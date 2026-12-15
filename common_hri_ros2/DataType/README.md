# DataType

## 概要

RoIS ComponentProfileで使用するデータ型を共通で管理するためのディレクトリである。

DataTypeList.xmlでは、各ComponentProfileのdata_type_refから参照されるデータ型について、識別ID、名称、分類およびデータ構造を定義する。

## ファイル構成

- DataTypeList.xml：データ型定義の一覧
- README.md：データ型定義の概要

## データ型の分類

- primitive：基本型
- enumeration：列挙型
- complex：複合型
- external：外部規格参照型
- set：集合型
- list：リスト型

## 定義方針

- データ型の名称、意味および構造はRoIS仕様書に基づく。
- データ型の識別IDは `urn:x-rois:def:DataType:rsdlab::` を使用する。
- ComponentProfileのdata_type_refとDataTypeListのidを対応付ける。
- 複数のコンポーネントで使用するデータ型は共通の定義を参照する。
- 外部規格で定義されるデータ型は、当該規格を参照する。

